"""Field overlays. All geometry uses metres, converted to the 1100-unit field."""
import math

from PyQt5.QtCore import QPointF, QRectF, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QPainter, QPen, QPolygonF, QPixmap, QTransform, QRegion
from PyQt5.QtWidgets import QWidget

from _field_paint_v4 import Overlay
from .field import paint_background, xy
from .placement import Placement


VERDICTS = {
    'inside': ('正确', '#007658', '#e1f5ed'),
    'overlap': ('越界', '#c3332e', '#ffebe7'),
    'outside': ('区外', '#b52938', '#ffe9ee'),
    'unknown': ('待判', '#966008', '#fff2cf'),
}
COLOR_LABEL = {'red': '红', 'blue': '蓝', 'mixed': '双色', 'unknown': '未知'}


def detail(o):
    layers = ' → '.join(COLOR_LABEL[c] for c in o['layers']) or '无法确定'
    margin = o['margin_m']
    edge = '无法估算' if margin is None else f'{margin*1000:+.1f} mm'
    return (f"#{o['id']:02d}  {o['name']}    {o['site'] or '—'}  "
            f"{VERDICTS[o['placement']][0]}\n自下而上  {layers}\n"
            f"估算边界余量  {edge}\n"
            f"X {o['x']:.3f}    Y {o['y']:.3f}    Z {o['z']:.3f} m\n"
            f"置信度 {o['confidence']:.0%}    已观测 {o['hits']} 次    {o['age']:.1f} 秒前")


class Map(QWidget):
    targetClicked = pyqtSignal(int)

    def __init__(self, field):
        super().__init__()
        self.field = field
        self.bg = None
        self.bg_size = None
        self.view_cache = None
        self._key = None
        self._bounds = QRectF()
        self._pulses = QRectF()
        self.sites = Placement(field).sites
        self.reserved = [QRectF(xy(s.x, s.y+s.size/2+.23).x()-31,
                                xy(s.x, s.y+s.size/2+.23).y()-13, 62, 26) for s in self.sites]
        self.overlay = Overlay([r.getRect() for r in self.reserved])
        self.setMinimumSize(400, 400)
        self.data = None
        self.selected = None
        self.connected = False
        self.setMouseTracking(True)
        self.hits = []

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            for rect, o in reversed(self.hits):
                if rect.contains(event.localPos()):
                    self.targetClicked.emit(o['id'])
                    return
            self.targetClicked.emit(-1)

    def mouseMoveEvent(self, event):
        point = event.localPos()
        target = next((o for rect, o in reversed(self.hits) if rect.contains(point)), None)
        self.setToolTip(detail(target) if target else '')

    def transform(self):
        side = min(self.width(), self.height())
        return QTransform().translate((self.width()-side)/2, (self.height()-side)/2).scale(
            side/1100, side/1100)

    def update_frame(self, data):
        previous = self.data if self.connected else None
        self.connected, self.data = True, data
        # Keep fresh hit-test metadata even when no visual field has changed.
        objects = data['objects']
        key = (self.selected, [(o['id'], o['kind'], o['name'], o['layers'], o['current'],
                               o['confirmed'], o['placement'], o['x'], o['y']) for o in objects])
        dirty = QRectF()
        if key != self._key:
            dirty = self._bounds
            self.layout_targets(objects)
            dirty = dirty.united(self._bounds)
            self._key = key
        else:
            latest = {o['id']: o for o in objects}
            self.hits = [(rect, latest[o['id']]) for rect, o in self.hits]
        pulse = QRectF()
        for event in reversed(data.get('events', [])):
            if data['stamp']-event['stamp'] > 2.5:
                break
            if event['action'] in ('removed', 'changed', 'picked'):
                pos = xy(event['x'], event['y'])
                pulse = pulse.united(QRectF(pos.x()-70, pos.y()-70, 140, 140))
        dirty = dirty.united(self._pulses).united(pulse)
        self._pulses = pulse
        if not previous or previous['state'] != data['state'] or previous['start'] != data['start']:
            self.update()
            return
        # In a moving scene both the old and the new footprints must be
        # repainted. The rest of the field stays in Qt's backing store.
        for key in ('view', 'trail'):
            if previous.get(key) != data.get(key):
                for source in (previous, data):
                    points = source.get(key)
                    if points:
                        box = QPolygonF([xy(*point) for point in points]).boundingRect()
                        dirty = dirty.united(box.adjusted(-6,-6,6,6))
        if previous['pose'][:4] != data['pose'][:4]:
            for source in (previous, data):
                pos = xy(*source['pose'][:2])
                dirty = dirty.united(QRectF(pos.x()-40, pos.y()-40, 80, 80))
        if not dirty.isEmpty():
            self.update(self.transform().mapRect(dirty).adjusted(-3,-3,3,3).toAlignedRect())

    def paintEvent(self, event):
        p = QPainter(self)
        transform = self.transform()
        ratio = self.devicePixelRatioF()
        size = (self.width(), self.height(), ratio)
        if self.bg_size != size:
            # Rasterise the static field at the actual display scale only on
            # resize or DPI changes. Discard the intermediate 1100-unit image.
            self.bg = QPixmap(round(self.width()*ratio), round(self.height()*ratio))
            self.bg.setDevicePixelRatio(ratio)
            self.bg.fill(Qt.transparent)
            painter = QPainter(self.bg)
            painter.setTransform(transform)
            painter.setRenderHints(QPainter.Antialiasing | QPainter.SmoothPixmapTransform)
            paint_background(painter, self.field)
            painter.end()
            self.bg_size = size
            self.view_cache = None
            self._key = None
        d = self.data
        view = d.get('view') if d and self.connected and d['state']=='running' else None
        # Reuse only the covered rectangle, never a second full-screen bitmap.
        if view and ratio == 1 and self.view_cache and self.view_cache[0] == view:
            if self.view_cache[1] is None:
                box = QPolygonF([xy(*point) for point in view]).boundingRect()
                rect = transform.mapRect(box).adjusted(-4,-4,4,4).toAlignedRect().intersected(self.rect())
                if not rect.isEmpty():
                    pix = self.bg.copy(rect)
                    layer = QPainter(pix)
                    layer.translate(-rect.x(), -rect.y())
                    layer.setTransform(transform, True)
                    layer.setRenderHints(QPainter.Antialiasing | QPainter.SmoothPixmapTransform)
                    self.draw_view(layer, view)
                    layer.end()
                    self.view_cache = (view, pix, rect)
        else:
            self.view_cache = (view, None)
        if self.view_cache[1] is None:
            p.drawPixmap(0, 0, self.bg)
        else:
            _, pix, rect = self.view_cache
            p.save()
            p.setClipRegion(QRegion(self.rect()).subtracted(QRegion(rect)))
            p.drawPixmap(0, 0, self.bg)
            p.restore()
            p.drawPixmap(rect.topLeft(), pix)
        p.setTransform(transform)
        p.setRenderHints(QPainter.Antialiasing | QPainter.SmoothPixmapTransform)
        if not d:
            return
        if self._key is None or self._key[0] != self.selected:
            self.layout_targets(d['objects'])
        if self.connected and d['state'] == 'running':
            if view and self.view_cache[1] is None:
                self.draw_view(p, view)
            self.draw_changes(p, d)
        if len(d['trail']) > 1:
            p.setPen(QPen(QColor('#137c85'), 4, Qt.DashLine))
            p.drawPolyline(QPolygonF([xy(*a) for a in d['trail']]))
        if not self.connected:
            p.setOpacity(.35)
        x, y, _, a = d['pose'][:4]
        if d['state'] in ('standby', 'calibrating'):
            x, y, _, deg = self.field['starts'][d['start']]
            a = math.radians(deg)
        self.draw_robot(p, xy(x, y), a, d['state'] == 'running')
        self.overlay.paint(p)

    @staticmethod
    def draw_view(p, points):
        if len(points) < 3:
            return
        p.save()
        p.setClipRect(QRectF(2, 2, 1096, 1096))
        p.setBrush(QColor(0, 174, 183, 39))
        p.setPen(QPen(QColor('#008996'), 3, Qt.DashLine, Qt.RoundCap, Qt.RoundJoin))
        p.drawPolygon(QPolygonF([xy(x, y) for x, y in points]))
        p.restore()

    @staticmethod
    def draw_changes(p, data):
        # A brief pulse marks a vanished footprint, never an inferred drop site.
        p.save()
        p.setClipRect(QRectF(2, 2, 1096, 1096))
        p.setBrush(Qt.NoBrush)
        for event in reversed(data.get('events', [])):
            age = data['stamp'] - event['stamp']
            if age > 2.5:
                break
            if event['action'] not in ('picked', 'removed', 'changed'):
                continue
            center = xy(event['x'], event['y'])
            radius = 34 + 12 * age
            p.setOpacity(max(0., min(1., 1.-age/2.5)))
            color = '#aa5b16' if event['action'] == 'removed' else '#165ca4'
            p.setPen(QPen(QColor(color), 4))
            p.drawEllipse(center, radius, radius)
        p.restore()

    @staticmethod
    def draw_robot(p, pos, yaw, running):
        p.save()
        p.translate(pos)
        p.rotate(-math.degrees(yaw))
        p.setPen(QPen(Qt.white, 4))
        p.setBrush(QColor('#00776c' if running else '#495d79'))
        p.drawPolygon(QPolygonF([QPointF(30, 0), QPointF(-22, -22),
                                 QPointF(-12, 0), QPointF(-22, 22)]))
        p.restore()

    def layout_targets(self, objects):
        hits, area = self.overlay.layout(objects, self.selected or -1, VERDICTS)
        transform = self.transform()
        self.hits = [(transform.mapRect(QRectF(x, y, 62, 60)), objects[i]) for i,x,y in hits]
        self._bounds = QRectF(*area)

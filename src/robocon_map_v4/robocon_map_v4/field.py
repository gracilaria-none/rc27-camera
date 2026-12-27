"""Static competition geometry. World +Y points north, screen +Y down."""
from mmap import mmap
from PyQt5 import sip
from .placement import Placement
from PyQt5.QtCore import QRectF, Qt, QPointF
from PyQt5.QtGui import QColor, QPen, QFont, QPainter, QPixmap, QImage


def xy(x, y):
    return QPointF(x * 100, (11-y)*100)


def box(x, y, w, h):
    return QRectF(x*100, (11-y-h)*100, w*100, h*100)


def label(p, x, y, text, size=19, color='#273c53'):
    p.setPen(QColor(color))
    f = QFont('Noto Sans CJK SC')
    f.setPixelSize(size)
    f.setWeight(QFont.DemiBold)
    p.setFont(f)
    p.drawText(box(x-1, y-.22, 2, .44), Qt.AlignCenter, text)


def paint_background(painter, field):
    # Use short-lived storage for the 4.6 MiB source raster. Consecutive
    # resizes otherwise leave a large spare allocation in the Qt process.
    with mmap(-1, 1100*1100*4) as pixels:
        # The unsized overload lets QImage draw into the supplied writable
        # buffer without detaching. Finish both paint operations before unmap.
        address = sip.voidptr(int(sip.voidptr(pixels)))
        image = QImage(address, 1100, 1100, 4400, QImage.Format_RGB32)
        background(field, image)
        painter.drawImage(0, 0, image)
        del image


def background(field, pix=None):
    if pix is None:
        pix = QPixmap(1100, 1100)
    pix.fill(Qt.white)
    p = QPainter(pix)
    p.setRenderHint(QPainter.Antialiasing)

    def rect(x, y, w, h, fill, edge=None):
        r = box(x, y, w, h)
        p.fillRect(r, QColor(fill))
        if edge:
            p.setPen(QPen(QColor(edge), 3))
            p.drawRect(r)

    for i, color in enumerate(('#fff3ef', '#edf5ff')):
        rect(i*5.5, 0, 5.5, 11, color)
    for x, y, side, z in field['platforms']:
        if z == .6:
            for i, color in enumerate(('#f9dcd7', '#d0e6fa')):
                rect(x+i*side/2, y, side/2, side, color)
        else:
            rect(x, y, side, side, '#eef2f6')
        p.setPen(QPen(QColor('#72859b'), 4))
        p.drawRect(box(x, y, side, side))

    for i, (x, c) in enumerate(((1.5, '#ffd496'), (8.5, '#add6fc'))):
        rect(i*9, 10, 2, 1, c)
        label(p, 1+i*9, 10.5, '储存区')
        rect(x, 4.7, 1, 3.5, ('#f3cbc2', '#b5d6fa')[i])
        rect(x, 3.7, 1, 1, c)
        label(p, x+.5, 6.45, '坡道')
        label(p, x+.5, 4.2, '传递区')
        for j in range(3):
            rect(x, 2.8+j*.3, 1, .3, ('#ffd6bd', '#a4daca')[i], '#ffffff')
        label(p, x+.5, 3.25, '阶梯')
    for y in (2.55, 7.7):
        rect(5, y, 1, .75, '#fff2cc')
    for lo, hi in ((0,.65),(1.85,2.5),(3.3,4),(7,7.7),(8.5,9.25),(10.25,11)):
        rect(5.485, lo, .03, hi-lo, '#6d7680')
    rect(4.9, .65, 1.2, 1.2, '#adb4b8')
    for i in range(5):
        for j in range(5):
            if (i+j)%2 == 0:
                rect(5+i*.2, .75+j*.2, .2, .2, '#334455' if i == j == 2 else '#fff4c7')
    rect(5, 9.25, 1, 1, '#bec4c6')
    for y in (9.75, 5.5):
        p.setPen(QPen(QColor('#624b31'), 4))
        p.setBrush(QColor('#ffce56'))
        p.drawEllipse(xy(5.5, y), 13.5, 13.5)
    p.setBrush(Qt.NoBrush)
    for i in range(1, 11):
        p.setPen(QPen(QColor(40, 57, 73, 24), 1, Qt.DashLine))
        p.drawLine(xy(i, 0), xy(i, 11))
        p.drawLine(xy(0, i), xy(11, i))
    for key, (x, y, _, _) in field['starts'].items():
        rect(x-.35, y-.35, .7, .7, '#ce4c51' if key[0]=='R' else '#386ab9')
        label(p, x, y, key, 22, '#ffffff')
    for site in Placement(field).sites:
        half = site.size / 2
        rect(site.x-half, site.y-half, site.size, site.size, '#b7ead4', '#228465')
        label(p, site.x, site.y+half+.23, site.name, 19, '#145844')
    for x,y,s in [(3.23,5.5,'L1'),(7.77,5.5,'L1'),(5.5,6.16,'L2'),
                  (6.1,10.65,'↑ 北'),(6.12,.32,'塔顶区'),(5.5,9,'五色石'),
                  (5.5,5.1,'中央基座'),(2.36,.35,'1 格 = 1 m')]:
        label(p,x,y,s,21)
    p.setPen(QPen(QColor('#475c71'), 5))
    p.drawRect(QRectF(0, 0, 1100, 1100))
    p.end()
    return pix

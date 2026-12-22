import json
import math
import sys
import signal
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from ament_index_python.packages import get_package_share_directory
from PyQt5.QtCore import Qt, QTimer, QPointF
from PyQt5.QtGui import QPainter, QPolygonF, QColor, QPen
from PyQt5.QtWidgets import (QApplication, QWidget, QLabel, QComboBox, QVBoxLayout,
                             QHBoxLayout, QPushButton, QTableWidget, QTableWidgetItem,
                             QHeaderView, QAbstractItemView)
from .field import background, xy, box, label
from .inputs import NAMES
from .mapper import config

STATES = dict(standby='待机',calibrating='静止校准',running='运行中',
              lost='定位中断',paused='暂停')


class Map(QWidget):
    def __init__(self,field):
        super().__init__()
        self.field = field
        self.bg = background(field)
        self.setMinimumSize(400,400)
        self.data = None

    def paintEvent(self,event):
        p = QPainter(self)
        side = min(self.width(),self.height())
        p.translate((self.width()-side)/2,(self.height()-side)/2)
        p.scale(side/1100,side/1100)
        p.setRenderHints(QPainter.Antialiasing|QPainter.SmoothPixmapTransform)
        p.drawPixmap(0,0,self.bg)
        d = self.data
        if not d:
            return
        p.setPen(QPen(QColor('#137c85'),4,Qt.DashLine))
        p.drawPolyline(QPolygonF([xy(*a) for a in d['trail']]))
        for o in d['objects']:
            x,y,k = o['x'],o['y'],int(o['code'])
            p.setOpacity(.48 if o['age']>.6 or not o['confirmed'] else 1.)
            w = .2 if k==3 else .35
            r = box(x-w/2,y-w/2,w,w)
            red,blue = QColor('#e03c42'),QColor('#195cf3')
            col = red if k in (1,23,24) else blue if k in (2,22,25) else QColor('#718096')
            p.fillRect(r,col)
            if k in (3,20,21):
                p.fillRect(box(x-w/2,y-w/2,w,w/2),red if k==21 else blue)
                p.fillRect(box(x-w/2,y,w,w/2),blue if k==21 else red)
            p.setPen(QPen(Qt.white,3))
            p.setBrush(Qt.NoBrush)
            p.drawRect(r)
            if k>=24:
                p.drawEllipse(xy(x,y),10,10)
            elif k>=20:
                p.drawLine(xy(x-w/2,y),xy(x+w/2,y))
            label(p,max(.25,min(x,10.75)),y+.33 if y<10.55 else y-.33,'#%d'%o['id'],22)
        p.setOpacity(1)
        x,y,_,a = d['pose'][:4]
        if d['state'] in ('standby','calibrating'):
            x,y,_,deg = self.field['starts'][d['start']]
            a = math.radians(deg)
        p.translate(xy(x,y))
        p.rotate(-math.degrees(a))
        p.setPen(QPen(QColor('#ffffff'),4))
        p.setBrush(QColor('#097574' if d['state']=='running' else '#465062'))
        p.drawPolygon(QPolygonF([QPointF(32,0),QPointF(-23,-22),QPointF(-12,0),QPointF(-23,22)]))


class Dashboard(QWidget):
    def __init__(self,node):
        super().__init__()
        path = Path(get_package_share_directory('robocon_map'))/'config/field.yaml'
        field = config(node.declare_parameter('field',str(path)).value)
        self.node = node
        self.pub = node.create_publisher(String,'/robocon_map/command',10)
        node.create_subscription(String,'/robocon_map/state',self.receive,1)
        self.last = 0
        self.setWindowTitle('ROBOCON 2027  ·  女娲补天')
        self.setStyleSheet('''
          QWidget { font: 14px "Noto Sans CJK SC"; background:#f3f6fa; color:#22364d; }
          QPushButton, QComboBox {padding:7px; border:1px solid #c7d3df; border-radius:5px; background:white;}
          QPushButton:hover {background:#dcf3ef;}
          QPushButton:disabled,QComboBox:disabled {color:#8a9bae; background:#ecf0f5;}
          QPushButton#go:enabled {background:#076c69;color:white;}
          QLabel#title {font-size:21px; font-weight:600;}
          QTableWidget {background:white; border:1px solid #d5dee7;}
          QHeaderView::section {background:#e0e8ef; padding:4px; border:none;}
        ''')
        main = QHBoxLayout(self)
        self.canvas = Map(field)
        main.addWidget(self.canvas,1)
        panel = QWidget()
        panel.setFixedWidth(366)
        main.addWidget(panel)
        controls = QVBoxLayout(panel)
        controls.setSpacing(9)
        title = QLabel('女娲补天   /   场地地图')
        title.setObjectName('title')
        controls.addWidget(title)
        self.status = QLabel('等待地图节点')
        self.position = QLabel('起点未确认')
        self.info = QLabel()
        self.warning = QLabel()
        self.warning.setWordWrap(True)
        self.warning.setStyleSheet('color:#a5490a')
        for w in (self.status,self.position,self.info,self.warning):
            controls.addWidget(w)
        self.selector = QComboBox()
        for key in field['starts']:
            self.selector.addItem(('红方' if key[0]=='R' else '蓝方')+' · '+key+
                                  ('  L1 重试' if key.endswith('3') else '  地面启动'),key)
        self.selector.activated.connect(lambda _:self.send('select '+self.selector.currentData()))
        controls.addWidget(self.selector)
        self.buttons = {}
        for group in [[('start','启动定位'),('pause','暂停'),('resume','恢复')],
                      [('retry','重试定位'),('clear','清除轨迹'),('reset','重置全场')]]:
            row = QHBoxLayout()
            for cmd,name in group:
                b = QPushButton(name)
                b.clicked.connect(lambda checked,k=cmd:self.send(k))
                self.buttons[cmd] = b
                row.addWidget(b)
            controls.addLayout(row)
        self.buttons['start'].setObjectName('go')
        self.sim = QWidget()
        buttons = QHBoxLayout(self.sim)
        buttons.setContentsMargins(0,0,0,0)
        for cmd,name in [('left','左转 45°'),('forward','前进 0.5 m'),('right','右转 45°')]:
            b = QPushButton(name)
            b.clicked.connect(lambda checked,k=cmd:self.send(k))
            buttons.addWidget(b)
        controls.addWidget(self.sim)
        controls.addWidget(QLabel('目标记录   ·   淡色表示历史或待确认'))
        self.table = QTableWidget(0,5)
        self.table.setHorizontalHeaderLabels(['编号','类别','X / m','Y / m','置信度'])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.verticalHeader().hide()
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setShowGrid(False)
        controls.addWidget(self.table,1)
        controls.addWidget(QLabel('▲ 机器人    ▪ 单箱    ⊟ 叠放    ⊙ 完整塔'))
        self.resize(1110,756)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.spin)
        self.timer.start(30)

    def send(self,cmd):
        self.pub.publish(String(data=cmd))

    def spin(self):
        if not rclpy.ok():
            self.close()
            return
        rclpy.spin_once(self.node,timeout_sec=0)
        if time.monotonic()-self.last>1:
            self.status.setText('地图节点未连接')
            self.warning.setText('等待数据，当前画面无效')

    def receive(self,msg):
        self.last = time.monotonic()
        d = self.canvas.data = json.loads(msg.data)
        self.canvas.update()
        st = d['state']
        sim = d['mode']=='sim'
        self.status.setText(('离线模拟' if sim else '实机')+'   /   '+STATES[st]+'   ·   '+d['source'])
        self.selector.setCurrentIndex(self.selector.findData(d['start']))
        self.selector.setEnabled(st in ('standby','paused','lost'))
        self.buttons['start'].setEnabled(st=='standby')
        self.buttons['pause'].setEnabled(st=='running')
        self.buttons['resume'].setEnabled(st=='paused')
        self.buttons['retry'].setEnabled(st in ('paused','lost','running'))
        self.sim.setVisible(sim)
        self.sim.setEnabled(st=='running' and not d['busy'])
        x,y,z,a,vx,vy = d['pose']
        self.position.setText(f'X {x:.2f}    Y {y:.2f} m    航向 {math.degrees(a):.1f}°    {math.hypot(vx,vy):.2f} m/s'
                              if st not in ('standby','calibrating') else '起点预览  ·  '+('静止就绪' if d['ready'] else '等待静止'))
        self.info.setText(f"IMU {d['hz']} Hz    观测 {d['fps']} Hz    丢弃 {d['dropped']} 帧")
        self.warning.setText(('位置可能漂移  ·  ' if d['warning'] else '')+d['message'])
        self.table.setRowCount(len(d['objects']))
        for i,o in enumerate(d['objects']):
            for j,value in enumerate(('%d'%o['id'],NAMES[int(o['code'])],f"{o['x']:.2f}",
                                      f"{o['y']:.2f}",f"{o['confidence']:.0%}")):
                item = self.table.item(i,j)
                if item is None:
                    item = QTableWidgetItem()
                    item.setTextAlignment(Qt.AlignCenter)
                    self.table.setItem(i,j,item)
                item.setText(value)
                item.setForeground(QColor('#738698' if o['age']>.6 or not o['confirmed'] else '#173651'))


def main():
    rclpy.init()
    app = QApplication(sys.argv)
    signal.signal(signal.SIGINT,lambda *_:app.quit())
    node = Node('field_dashboard')
    ui = Dashboard(node)
    ui.show()
    try:
        app.exec_()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

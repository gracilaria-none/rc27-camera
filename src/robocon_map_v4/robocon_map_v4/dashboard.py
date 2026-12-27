"""ROS 2 monitor for field projections and placement estimates."""
import json
import math
from pathlib import Path
import signal
import sys
import time
import yaml

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, String
from ament_index_python.packages import get_package_share_directory
from PyQt5.QtCore import Qt, QTimer, QEvent
from PyQt5.QtGui import QColor
from PyQt5.QtWidgets import (
    QApplication, QAbstractItemView, QComboBox, QFrame, QHBoxLayout, QHeaderView,
    QLabel, QPushButton, QSizePolicy, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget, QToolTip,
)

from .canvas import Map, VERDICTS, COLOR_LABEL, detail

STATES = dict(standby='待机', calibrating='静止校准', running='运行中',
              lost='定位中断', paused='暂停')
GRASP = {
    'UNKNOWN': ('待确认', '#526780', '#edf2f8'),
    'GRASPED': ('已抓住', '#006d51', '#daf6e9'),
    'NOT_GRASPED': ('未抓住', '#a25d06', '#fff1d0'),
    'DROPPED': ('掉落待确认', '#b32938', '#ffe9ee'),
}
STYLE = """
QWidget { font: 14px "Noto Sans CJK SC"; color:#223951; }
QWidget#dashboard { background:#edf2f7; }
QFrame#panel { background:white; border:1px solid #dbe3ec; border-radius:12px; }
QFrame#header { background:#142b44; }
QLabel#title { color:white; font-size:21px; font-weight:700; }
QLabel#sub { color:#b6cee5; font-size:14px; }
QLabel#status { background:#23425c; color:white; font-weight:600; padding:6px 12px; border-radius:6px; }
QLabel#section { font-size:16px; font-weight:700; color:#112c46; }
QLabel#muted { color:#526a83; font-size:13px; }
QLabel#message { color:#10735f; font-size:13px; }
QComboBox, QPushButton { padding:4px 6px; border:1px solid #cfdce6; border-radius:6px; background:white; }
QPushButton:hover, QComboBox:hover { background:#e1f4f4; border-color:#82b9b9; }
QPushButton:pressed { background:#cce6ea; }
QPushButton:disabled, QComboBox:disabled {color:#8899ab; background:#f3f6f9; border-color:#e2e9f0;}
QComboBox QAbstractItemView { background:white; selection-background-color:#d8edff; selection-color:#152941; }
QPushButton#go:enabled {background:#007965; color:white; font-weight:600; border-color:#007965;}
QPushButton#go:hover:enabled { background:#006451; }
QPushButton#demo:enabled {color:#0e5a94; background:#eaf4ff; border-color:#b2d6f4; font-weight:600; }
QPushButton#demo:hover:enabled {background:#d9ecff;}
QPushButton#target:enabled {background:#165ca4; color:white; border-color:#165ca4; font-weight:600;}
QPushButton#target:hover:enabled { background:#134b83; }
QTableWidget {background:white; alternate-background-color:#f6f9fc; border:none; selection-background-color:#d4ecfa; selection-color:#163d5a;}
QHeaderView::section {background:#edf2f7; color:#475d76; padding:5px 0px; font-size:13px; font-weight:600; border:none;}
QTableWidget::item {padding:0px; border:none;}
QToolTip {background:#132c44; color:white; padding:6px; border:none;}
"""


def label(text='', style='muted'):
    widget = QLabel(text)
    widget.setObjectName(style)
    return widget


def panel(parent, margin=10):
    frame = QFrame()
    frame.setObjectName('panel')
    layout = QVBoxLayout(frame)
    layout.setContentsMargins(margin, margin, margin, margin)
    layout.setSpacing(6)
    parent.addWidget(frame)
    return layout


def row(parent, *widgets):
    layout = QHBoxLayout()
    layout.setSpacing(8)
    for widget in widgets:
        if widget is None:
            layout.addStretch()
        else:
            layout.addWidget(widget)
    parent.addLayout(layout)
    return layout


def flexible_label(text='', style='muted'):
    widget = label(text, style)
    widget.setTextFormat(Qt.PlainText)
    widget.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
    return widget


def recency(age):
    if age < 1:
        return '刚刚'
    if age < 60:
        return f'{int(age)} 秒前'
    if age < 3600:
        return f'{int(age//60)} 分前'
    return f'{int(age//3600)} 时前'


class TargetTable(QTableWidget):
    """Resolve hover details from the latest message without repainting seven cells."""
    objects = ()

    def viewportEvent(self, event):
        if event.type() == QEvent.ToolTip:
            row = self.indexAt(event.pos()).row()
            if 0 <= row < len(self.objects):
                QToolTip.showText(event.globalPos(), detail(self.objects[row]), self.viewport())
                return True
        return super().viewportEvent(event)


class Dashboard(QWidget):
    def __init__(self, node):
        super().__init__()
        path = Path(get_package_share_directory('robocon_map_v4'))/'config/field.yaml'
        field = yaml.safe_load(Path(node.declare_parameter('field', str(path)).value).read_text())
        topic = '/' + node.declare_parameter('map_node', 'robocon_map_v3').value
        self.node = node
        self.pub = node.create_publisher(String, topic + '/command', 10)
        self.grasp_target = node.create_publisher(Int32, topic + '/grasp_target', 10)
        node.create_subscription(String, topic + '/state', self.receive, 1)
        self.last = 0.
        self.setObjectName('dashboard')
        self.setWindowTitle('ROBOCON 2027 · 女娲补天 | 建塔区域监测 V4')
        self.setStyleSheet(STYLE)
        self.buttons = {}
        self.counters = {}
        main = QVBoxLayout(self)
        main.setContentsMargins(0, 0, 0, 0)
        main.setSpacing(0)
        header = QFrame()
        header.setObjectName('header')
        bar = QHBoxLayout(header)
        bar.setContentsMargins(20, 10, 20, 10)
        bar.setSpacing(18)
        bar.addWidget(label('女娲补天  /  场地地图', 'title'))
        bar.addWidget(label('ROBOCON 2027    ·    V4', 'sub'))
        bar.addStretch()
        self.info = label('', 'sub')
        self.status = label('等待地图节点', 'status')
        bar.addWidget(self.info)
        bar.addWidget(self.status)
        main.addWidget(header)
        body = QHBoxLayout()
        body.setContentsMargins(14, 14, 14, 14)
        body.setSpacing(14)
        main.addLayout(body, 1)
        left = panel(body, 12)
        body.setStretch(0, 1)
        self.scene = label('等待数据')
        row(left, label('赛场俯视图', 'section'), self.scene, None,
            label('绿色方框为建塔处   ·   单位 m'))
        self.canvas = Map(field)
        left.addWidget(self.canvas, 1)
        self.view_label = label('暂无视野', 'message')
        row(left, label('▲ 机器人   ·   图层自下而上   ·   灰色层为未知色'), None, self.view_label)
        right = QVBoxLayout()
        right.setSpacing(9)
        body.addLayout(right)
        summary = panel(right)
        self.total = label('当前 0 个目标')
        row(summary, label('区域判定', 'section'), self.total, None, label('仅统计已确认目标   ·   投影估算'))
        counts = QHBoxLayout()
        counts.setSpacing(8)
        summary.addLayout(counts)
        for status, (name, ink, bg) in VERDICTS.items():
            card = QLabel()
            card.setAlignment(Qt.AlignCenter)
            card.setStyleSheet(f'background:{bg};color:{ink};border-radius:7px;padding:4px 2px;')
            counts.addWidget(card, 1)
            self.counters[status] = card
        self.set_counts({})
        self.event = flexible_label('等待观测')
        row(summary, label('地图动态', 'message'), self.event).setStretch(1, 1)
        records = panel(right)
        right.setStretch(1, 1)
        row(records, label('目标记录', 'section'), None, label('点击行定位   ·   淡色为历史或待确认'))
        self.rows = []
        self.table = TargetTable(0, 7)
        self.table.setHorizontalHeaderLabels(['编号', '类型', '建塔处', '判定', 'X / Y (m)', '置信度', '最近观测'])
        self.table.verticalHeader().hide()
        self.table.verticalHeader().setMinimumSectionSize(25)
        self.table.verticalHeader().setDefaultSectionSize(27)
        self.table.horizontalHeader().setMinimumSectionSize(36)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Fixed)
        for j, width in enumerate((43, 82, 59, 54, 102, 54, 72)):
            self.table.setColumnWidth(j, width)
        self.table.horizontalHeader().setSectionResizeMode(4, QHeaderView.Stretch)
        self.table.setMinimumWidth(489)
        self.table.setAlternatingRowColors(True)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.table.setShowGrid(False)
        self.table.itemSelectionChanged.connect(self.highlight)
        self.canvas.targetClicked.connect(self.select_target)
        records.addWidget(self.table, 1)
        self.inspector = label()
        records.addWidget(self.inspector)
        self.empty = QLabel('暂无目标', self.table.viewport())
        self.empty.setAlignment(Qt.AlignCenter)
        self.empty.setObjectName('muted')
        self.empty.setAttribute(Qt.WA_TransparentForMouseEvents)
        grasp = panel(right)
        self.grasp_status = label('待确认')
        self.grasp_item = flexible_label('未指定目标')
        self.grasp_message = flexible_label('选择目标，点击「指定抓取」关联抓取反馈。')
        target = self.button('target', '指定抓取')
        target.setObjectName('target')
        target.setToolTip('将选中目标的地图编号发送给地图节点，不控制机械臂。')
        row(grasp, label('抓取反馈', 'section'), self.grasp_status,
            self.grasp_item, target).setStretch(2, 1)
        grasp.addWidget(self.grasp_message)
        self.test_grasp = QWidget()
        sim_buttons = QHBoxLayout(self.test_grasp)
        sim_buttons.setContentsMargins(0, 0, 0, 0)
        for cmd, name in [('pick', '模拟抓住'), ('miss', '模拟空抓'),
                          ('drop', '模拟掉落'), ('change', '场地变化')]:
            sim_buttons.addWidget(self.button(cmd, name))
        grasp.addWidget(self.test_grasp)
        self.grasp_panel = grasp.parentWidget()
        self.grasp_panel.setEnabled(False)
        controls = panel(right)
        self.warning = flexible_label('等待定位数据', 'message')
        self.warning.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        row(controls, label('定位与控制', 'section'), self.warning).setStretch(1, 1)
        self.position = label('起点未确认')
        controls.addWidget(self.position)
        self.selector = QComboBox()
        for key in field['starts']:
            self.selector.addItem(('红方' if key[0] == 'R' else '蓝方') + '  ·  ' + key +
                                  ('   L1 重试' if key.endswith('3') else '   地面启动'), key)
        self.selector.activated.connect(lambda _: self.send('select '+self.selector.currentData()))
        row(controls, self.selector, self.button('start', '启动定位'),
            self.button('pause', '暂停'), self.button('resume', '恢复'))
        self.buttons['start'].setObjectName('go')
        row(controls, self.button('retry', '重试定位'), self.button('clear', '清除轨迹'),
            self.button('reset', '重置全场'))
        self.sim = QWidget()
        buttons = QHBoxLayout(self.sim)
        buttons.setContentsMargins(0, 0, 0, 0)
        for cmd, name in [('left', '左转 45°'), ('forward', '前进 0.5 m'),
                          ('right', '右转 45°'), ('demo', '区域示例')]:
            buttons.addWidget(self.button(cmd, name))
        self.buttons['demo'].setObjectName('demo')
        controls.addWidget(self.sim)
        self.controls = controls.parentWidget()
        self.controls.setEnabled(False)
        self.test_grasp.hide()
        self.sim.hide()
        self.sections = (summary, records, grasp, controls)
        self.compact = None
        screen = QApplication.primaryScreen().availableGeometry()
        self.resize(min(1336, screen.width()-32), min(900, screen.height()-64))
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.spin)
        self.timer.start(30)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        compact = self.height() < 800
        if compact == self.compact:
            return
        self.compact = compact
        margin = 6 if compact else 10
        for section in self.sections:
            section.setContentsMargins(margin, margin, margin, margin)
            section.setSpacing(3 if compact else 6)
        self.table.verticalHeader().setDefaultSectionSize(25 if compact else 27)

    def button(self, cmd, name):
        button = QPushButton(name)
        button.clicked.connect(lambda checked, k=cmd: self.send(k))
        self.buttons[cmd] = button
        return button

    def set_counts(self, values):
        self.total.setText(f'当前 {sum(values.values())} 个目标')
        for key, widget in self.counters.items():
            widget.setText(f'{VERDICTS[key][0]} &nbsp;'
                           f'<span style="font-size:21px;font-weight:700">{values.get(key, 0)}</span>')

    def select_target(self, ident):
        for i in range(self.table.rowCount()):
            if self.table.item(i, 0).data(Qt.UserRole) == ident:
                self.table.selectRow(i)
                self.table.scrollToItem(self.table.item(i, 0))
                return
        self.table.clearSelection()

    def highlight(self):
        selected = self.table.selectedItems()
        self.canvas.selected = selected[0].data(Qt.UserRole) if selected else None
        self.canvas._key = None
        self.canvas.update()
        self.update_inspector()

    def update_inspector(self):
        objects = self.canvas.data['objects'] if self.canvas.data else ()
        target = next((o for o in objects if o['id'] == self.canvas.selected), None)
        d = self.canvas.data or {}
        ready = self.canvas.connected and d.get('state') == 'running'
        available = bool(ready and target and target['current'] and target['kind'] != 'unknown')
        self.buttons['target'].setEnabled(available)
        sim = ready and d.get('mode') == 'sim' and not d.get('busy')
        held = d.get('grasp', {}).get('held', False)
        self.buttons['pick'].setEnabled(sim and available)
        self.buttons['miss'].setEnabled(sim and available)
        self.buttons['drop'].setEnabled(sim and held)
        self.buttons['change'].setEnabled(sim)
        if target is None:
            self.inspector.setText('选择图标或记录，查看各层颜色与边界余量。')
            return
        colors = ' → '.join(COLOR_LABEL[c] for c in target['layers']) or '未知'
        m = target['margin_m']
        edge = '无法估算' if m is None else f'{1000*m:+.1f} mm'
        self.inspector.setText(f"#{target['id']:02d}    自下而上  {colors}     ·     边界余量  {edge}")

    def send(self, cmd):
        if not self.canvas.connected:
            return
        if cmd in ('pick', 'miss', 'drop', 'change') and self.canvas.data['mode'] != 'sim':
            return
        if cmd in ('target', 'pick', 'miss'):
            ident = self.canvas.selected
            if not any(o['id'] == ident and o['current'] and o['kind'] != 'unknown'
                       for o in self.canvas.data['objects']):
                return
            if cmd == 'target':
                self.grasp_target.publish(Int32(data=ident))
                return
            cmd += f' {ident}'
        self.pub.publish(String(data=cmd))

    def show_feedback(self, d, previous=None):
        # The event ages still change when the grasp state stays the same.
        if (not previous or d.get('grasp') != previous.get('grasp')
                or d.get('showcase') != previous.get('showcase')
                or bool(d.get('view')) != bool(previous.get('view'))):
            self.show_grasp(d)
        events = d.get('events', [])
        lines = [f"{recency(max(0., d['stamp'] - e['stamp']))}    {e['message']}"
                 for e in reversed(events[-8:])]
        self.event.setText(lines[0] if lines else '暂无变化')
        self.event.setToolTip('\n'.join(lines))

    def show_grasp(self, d):
        grasp = d.get('grasp', {})
        state = 'DROPPED' if grasp.get('drop_pending') else grasp.get('status', 'UNKNOWN')
        name, ink, bg = GRASP.get(state, GRASP['UNKNOWN'])
        if self.grasp_status.text() != name or not self.grasp_status.styleSheet():
            self.grasp_status.setText(name)
            self.grasp_status.setStyleSheet(
                f'color:{ink};background:{bg};border-radius:5px;font-weight:600;padding:3px 7px;')
        ident = grasp.get('target_id')
        target = f'#{ident:02d}' if ident else '未指定目标'
        item = grasp.get('item', '')
        self.grasp_item.setText(f'{target}    {item}')
        self.grasp_item.setToolTip(self.grasp_item.text())
        self.grasp_message.setText(grasp.get('message') or '选择目标，点击「指定抓取」关联抓取反馈。')
        self.grasp_message.setToolTip(self.grasp_message.text())
        self.view_label.setText('多视角区域示例' if d.get('showcase') else
                                '青色覆盖为相机视野' if d.get('view') else '暂无视野')

    def spin(self):
        if not rclpy.ok():
            self.close()
            return
        rclpy.spin_once(self.node, timeout_sec=0)
        if time.monotonic()-self.last > 1 and self.canvas.connected:
            self.status.setText('地图节点未连接')
            self.warning.setText('等待数据，当前画面无效')
            self.info.clear()
            self.set_counts({})
            self.controls.setEnabled(False)
            self.grasp_panel.setEnabled(False)
            self.grasp_status.setText('未连接')
            self.grasp_status.setStyleSheet('')
            self.grasp_item.clear()
            self.grasp_message.setText('抓取反馈已失效')
            self.view_label.setText('暂无视野')
            self.event.setText('等待地图节点连接')
            self.canvas.connected = False
            self.canvas.update()
            self.table.setEnabled(False)

    def receive(self, msg):
        self.last = time.monotonic()
        d = json.loads(msg.data)
        previous = self.canvas.data
        reconnect = not self.canvas.connected
        if (not self.canvas.connected or d['state'] == 'standby' or
                previous and previous['showcase'] != d['showcase']):
            self.table.clearSelection()
        self.canvas.update_frame(d)
        st = d['state']
        sim = d['mode'] == 'sim'
        if reconnect or not previous or any(d[k] != previous[k] for k in
                                            ('state','start','mode','showcase','source')):
            self.controls.setEnabled(True)
            self.grasp_panel.setEnabled(True)
            self.table.setEnabled(True)
            self.status.setText(('模拟' if sim else '实机')+'  ·  '+STATES[st])
            scene = '区域示例' if d['showcase'] else ('随车模拟' if sim else '实机观测')
            self.scene.setText(scene+'   /   '+('三维检测' if d['source']=='detections' else '目标矩阵'))
            self.selector.setCurrentIndex(self.selector.findData(d['start']))
            self.selector.setEnabled(st in ('standby', 'paused', 'lost'))
            self.buttons['start'].setEnabled(st == 'standby')
            self.buttons['pause'].setEnabled(st == 'running')
            self.buttons['resume'].setEnabled(st == 'paused')
            self.buttons['retry'].setEnabled(st in ('paused', 'lost', 'running'))
            self.buttons['demo'].setText('随车模拟' if d['showcase'] else '区域示例')
            self.sim.setVisible(sim)
            self.test_grasp.setVisible(sim)
        self.sim.setEnabled(st == 'running' and not d['busy'])
        x, y, z, a, vx, vy = d['pose']
        self.position.setText(f'X  {x:.2f} m      Y  {y:.2f} m      航向  {math.degrees(a):.1f}°      速度  {math.hypot(vx,vy):.2f} m/s'
                              if st not in ('standby', 'calibrating') else '起点预览  ·  '+('静止就绪' if d['ready'] else '等待静止'))
        self.info.setText(f"IMU  {d['hz']} Hz      观测  {d['fps']} Hz      丢弃  {d['dropped']} 帧")
        self.warning.setText(('位置可能漂移  ·  ' if d['warning'] else '')+d['message'])
        self.warning.setToolTip(self.warning.text())
        style = 'color:#a5490a' if d['warning'] or st=='lost' else ''
        if style != self.warning.styleSheet():
            self.warning.setStyleSheet(style)
        if previous is None or previous['counts'] != d['counts'] or reconnect:
            self.set_counts(d['counts'])
        self.show_feedback(d, None if reconnect else previous)
        self.fill_table(d['objects'])
        self.update_inspector()

    def fill_table(self, objects):
        self.empty.setGeometry(self.table.viewport().rect())
        self.empty.setVisible(not objects)
        self.table.objects = objects
        if len(objects) != self.table.rowCount():
            self.table.setRowCount(len(objects))
        rows = []
        for i, o in enumerate(objects):
            status, ink, bg = VERDICTS[o['placement']]
            region = o['site'] or '—'
            text = (f"#{o['id']:02d}", o['name'], region, status,
                    f"{o['x']:.2f} / {o['y']:.2f}", f"{o['confidence']:.0%}", recency(o['age']))
            signature = (text, o['id'], o['current'])
            rows.append(signature)
            prev = self.rows[i] if i < len(self.rows) else None
            if prev == signature:
                continue
            for j, value in enumerate(text):
                if prev and prev[1:] == signature[1:] and prev[0][j] == value:
                    continue
                item = self.table.item(i, j)
                if item is None:
                    item = QTableWidgetItem()
                    item.setTextAlignment(Qt.AlignCenter)
                    self.table.setItem(i, j, item)
                if not prev or prev[1] != o['id']:
                    item.setData(Qt.UserRole, o['id'])
                item.setText(value)
                if not prev or prev[2] != o['current'] or j == 3:
                    color = ink if j == 3 else '#203951'
                    item.setForeground(QColor(color if o['current'] else '#8997a7'))
                    if j == 3:
                        item.setBackground(QColor(bg if o['current'] else '#edf1f5'))
        self.rows = rows
        if self.canvas.selected is not None:
            selected = self.table.selectedItems()
            if not selected or selected[0].data(Qt.UserRole) != self.canvas.selected:
                self.select_target(self.canvas.selected)


def main():
    rclpy.init()
    app = QApplication(sys.argv)
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    node = Node('field_dashboard_v4')
    ui = Dashboard(node)
    ui.show()
    try:
        app.exec_()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

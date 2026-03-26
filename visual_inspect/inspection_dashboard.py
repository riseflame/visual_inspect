"""
PyQt5 可视化检测控制仪表盘

提供以下功能:
  - 模型位姿调整 (XYZ + RPY)
  - Plan / Execute / Home 操作按钮
  - 视点可达性状态表格 (灰色=待定, 绿色=可达, 红色=不可达/失败, 橙色=执行中, 蓝色=已执行)
  - 实时操作日志

线程架构:
  - ROS2 节点在后台线程中 spin
  - Qt 事件循环在主线程中运行
  - 通过 RosBridge (pyqtSignal) 实现跨线程安全通信
"""

import json
import signal
import sys
import threading

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import PoseStamped, PoseArray
from std_msgs.msg import Int32, String
from std_srvs.srv import Trigger

from PyQt5.QtCore import Qt, QTimer, pyqtSignal, QObject
from PyQt5.QtGui import QFont, QColor
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QGroupBox, QLabel, QPushButton, QDoubleSpinBox, QTableWidget,
    QTableWidgetItem, QTextEdit, QSplitter, QHeaderView, QGridLayout,
    QProgressBar, QFrame,
)

from visual_inspect.viewpoint_utils import (
    load_viewpoints, rotation_matrix_to_quaternion, quaternion_to_rotation_matrix,
)


# --------------------------------------------------------------------------
# 线程安全桥接: ROS2 回调线程 → Qt 主线程
# ROS2 回调在 MultiThreadedExecutor 的工作线程中触发,
# 不能直接操作 Qt 控件. pyqtSignal 自动跨线程投递.
# --------------------------------------------------------------------------
class RosBridge(QObject):
    """将 ROS2 回调中的数据通过 Qt 信号安全传递到 GUI 线程."""
    log_signal = pyqtSignal(str)
    targets_signal = pyqtSignal(int)         # 接收到的目标位姿数量
    plan_result_signal = pyqtSignal(str)     # 规划服务响应 (JSON 字符串)
    exec_result_signal = pyqtSignal(str)     # 单视点执行结果 (JSON)


class DashboardNode(Node):
    """ROS2 节点: 发布模型位姿, 调用规划服务, 发送执行命令, 接收结果."""
    def __init__(self, bridge: RosBridge):
        super().__init__('inspection_dashboard')
        self.bridge = bridge
        self._cb = ReentrantCallbackGroup()

        self.create_subscription(
            PoseArray, '/camera_target_poses', self._targets_cb, 10)

        self.pose_pub = self.create_publisher(PoseStamped, '/model_pose', 10)

        self._plan_cli = self.create_client(
            Trigger, '/plan_inspection', callback_group=self._cb)
        self._vp_cmd_pub = self.create_publisher(
            Int32, '/execute_viewpoint_cmd', 10)
        self.create_subscription(
            String, '/execute_viewpoint_result', self._vp_result_cb, 10)

    def publish_model_pose(self, x, y, z, roll, pitch, yaw):
        """RPY 转四元数并发布 /model_pose, 驱动 planner 和 visualizer 更新."""
        cr, sr = np.cos(roll), np.sin(roll)
        cp, sp = np.cos(pitch), np.sin(pitch)
        cy, sy = np.cos(yaw), np.sin(yaw)
        R = np.array([
            [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
            [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
            [-sp,   cp*sr,            cp*cr],
        ])
        q = rotation_matrix_to_quaternion(R)

        msg = PoseStamped()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.position.z = z
        msg.pose.orientation.x = float(q[0])
        msg.pose.orientation.y = float(q[1])
        msg.pose.orientation.z = float(q[2])
        msg.pose.orientation.w = float(q[3])
        self.pose_pub.publish(msg)

    def call_plan(self):
        if not self._plan_cli.wait_for_service(timeout_sec=2.0):
            self.bridge.plan_result_signal.emit('Service /plan_inspection not available')
            return
        future = self._plan_cli.call_async(Trigger.Request())
        future.add_done_callback(self._plan_done)

    def execute_single_vp(self, index: int):
        msg = Int32()
        msg.data = index
        self._vp_cmd_pub.publish(msg)

    def _plan_done(self, future):
        try:
            resp = future.result()
            self.bridge.plan_result_signal.emit(resp.message)
        except Exception as e:
            self.bridge.plan_result_signal.emit(f'Error: {e}')

    def _vp_result_cb(self, msg):
        self.bridge.exec_result_signal.emit(msg.data)

    def _targets_cb(self, msg):
        self.bridge.targets_signal.emit(len(msg.poses))


# --------------------------------------------------------------------------
# Main window
# --------------------------------------------------------------------------
class DashboardWindow(QMainWindow):
    def __init__(self, node: DashboardNode, bridge: RosBridge,
                 viewpoints: list):
        super().__init__()
        self.node = node
        self.bridge = bridge
        self.viewpoints = viewpoints
        self.setWindowTitle('Visual Inspection Dashboard')
        self.setMinimumSize(480, 680)

        self._vp_reachable = [False] * len(viewpoints)  # 各视点可达性标志
        self._planned = False  # 是否已完成规划

        self._build_ui()
        self._connect_signals()

        # 5Hz 定时发布 /model_pose, 使 model_visualizer 能持续广播 TF
        self._pose_timer = QTimer(self)
        self._pose_timer.timeout.connect(self._publish_pose)
        self._pose_timer.start(200)  # 200ms = 5 Hz

    # ------------------------------------------------------------------
    def _build_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        layout = QVBoxLayout(central)
        layout.setSpacing(8)

        # ── Title ─────────────────────────────────────────────────
        title = QLabel('Visual Inspection Control')
        title.setFont(QFont('Sans', 14, QFont.Bold))
        title.setAlignment(Qt.AlignCenter)
        layout.addWidget(title)

        # ── Model Pose ────────────────────────────────────────────
        pose_group = QGroupBox('Model Position')
        pg = QGridLayout(pose_group)

        labels = ['X (m)', 'Y (m)', 'Z (m)', 'Roll (°)', 'Pitch (°)', 'Yaw (°)']
        defaults = [0.0, 0.18, 0.065, 0.0, 0.0, 0.0]
        ranges = [(-1, 1), (-1, 1), (-0.5, 1), (-180, 180), (-180, 180), (-180, 180)]
        self.pose_spins = []

        for i, (lbl, default, (lo, hi)) in enumerate(zip(labels, defaults, ranges)):
            col = (i % 3) * 2
            row = i // 3
            pg.addWidget(QLabel(lbl), row, col)
            spin = QDoubleSpinBox()
            spin.setRange(lo, hi)
            spin.setSingleStep(0.01 if i < 3 else 5.0)
            spin.setDecimals(4 if i < 3 else 1)
            spin.setValue(default)
            spin.valueChanged.connect(self._publish_pose)
            pg.addWidget(spin, row, col + 1)
            self.pose_spins.append(spin)

        layout.addWidget(pose_group)

        # ── Action Buttons ────────────────────────────────────────
        btn_layout = QHBoxLayout()

        self.btn_plan = QPushButton('Plan Inspection')
        self.btn_plan.setStyleSheet(
            'QPushButton{background:#4CAF50;color:white;padding:10px;'
            'font-weight:bold;border-radius:4px}'
            'QPushButton:hover{background:#45a049}'
            'QPushButton:disabled{background:#888}')
        btn_layout.addWidget(self.btn_plan)

        self.btn_exec = QPushButton('Execute Selected')
        self.btn_exec.setEnabled(False)
        self.btn_exec.setStyleSheet(
            'QPushButton{background:#2196F3;color:white;padding:10px;'
            'font-weight:bold;border-radius:4px}'
            'QPushButton:hover{background:#1e88e5}'
            'QPushButton:disabled{background:#888}')
        btn_layout.addWidget(self.btn_exec)

        self.btn_stop = QPushButton('Home')
        self.btn_stop.setStyleSheet(
            'QPushButton{background:#FF9800;color:white;padding:10px;'
            'font-weight:bold;border-radius:4px}'
            'QPushButton:hover{background:#fb8c00}')
        btn_layout.addWidget(self.btn_stop)

        layout.addLayout(btn_layout)

        # ── Progress ──────────────────────────────────────────────
        self.progress = QProgressBar()
        self.progress.setTextVisible(True)
        self.progress.setFormat('Idle')
        self.progress.setValue(0)
        layout.addWidget(self.progress)

        # ── Viewpoint Table ───────────────────────────────────────
        vp_group = QGroupBox(f'Viewpoints ({len(self.viewpoints)})')
        vg = QVBoxLayout(vp_group)

        self.table = QTableWidget(len(self.viewpoints), 4)
        self.table.setHorizontalHeaderLabels(['ID', 'Region', 'Points', 'Status'])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.table.setSelectionBehavior(QTableWidget.SelectRows)
        self.table.setSelectionMode(QTableWidget.SingleSelection)
        self.table.setAlternatingRowColors(True)
        self.table.verticalHeader().setVisible(False)

        for row, vp in enumerate(self.viewpoints):
            self.table.setItem(row, 0, QTableWidgetItem(str(vp['id'])))
            self.table.setItem(row, 1, QTableWidgetItem(str(vp['region_id'])))
            self.table.setItem(row, 2, QTableWidgetItem(str(vp['n_points'])))
            status = QTableWidgetItem('Pending')
            status.setForeground(QColor('#999'))
            self.table.setItem(row, 3, status)

        vg.addWidget(self.table)
        layout.addWidget(vp_group)

        # ── Log ───────────────────────────────────────────────────
        log_group = QGroupBox('Log')
        lg = QVBoxLayout(log_group)
        self.log_text = QTextEdit()
        self.log_text.setReadOnly(True)
        self.log_text.setMaximumHeight(120)
        self.log_text.setFont(QFont('Monospace', 9))
        lg.addWidget(self.log_text)
        layout.addWidget(log_group)

    # ------------------------------------------------------------------
    def _connect_signals(self):
        self.btn_plan.clicked.connect(self._on_plan)
        self.btn_exec.clicked.connect(self._on_exec)
        self.btn_stop.clicked.connect(self._on_home)

        self.bridge.plan_result_signal.connect(self._on_plan_result)
        self.bridge.exec_result_signal.connect(self._on_exec_result)
        self.bridge.targets_signal.connect(self._on_targets)
        self.bridge.log_signal.connect(self._log)

        self.table.itemSelectionChanged.connect(self._on_selection_changed)

    # ------------------------------------------------------------------
    def _publish_pose(self):
        if not rclpy.ok():
            self._pose_timer.stop()
            return
        vals = [s.value() for s in self.pose_spins]
        self.node.publish_model_pose(
            vals[0], vals[1], vals[2],
            np.radians(vals[3]), np.radians(vals[4]), np.radians(vals[5]))

    def _on_plan(self):
        self.btn_plan.setEnabled(False)
        self.btn_exec.setEnabled(False)
        self._planned = False
        self.progress.setFormat('Planning...')
        self.progress.setValue(0)
        self._reset_table_status()
        self._log('Sending plan request...')
        threading.Thread(target=self.node.call_plan, daemon=True).start()

    def _on_exec(self):
        rows = self.table.selectionModel().selectedRows()
        if not rows:
            self._log('Please select a viewpoint row first')
            return
        row = rows[0].row()
        if not self._vp_reachable[row]:
            self._log(f'VP {self.viewpoints[row]["id"]} is not reachable')
            return
        self.btn_exec.setEnabled(False)
        self.btn_plan.setEnabled(False)
        self._set_vp_status(row, 'Executing...', '#FF9800')
        self.progress.setFormat(f'Executing VP {self.viewpoints[row]["id"]}...')
        self._log(f'Executing VP {self.viewpoints[row]["id"]}...')
        self.node.execute_single_vp(row)

    def _on_home(self):
        self._log('Requesting home position...')
        # Call plan service as a way to reset, or publish a dedicated topic
        # For now, exec will return home at the end; just log intent
        self._log('Home command: re-launch or call /execute_inspection which returns to init.')

    def _on_plan_result(self, message: str):
        self.btn_plan.setEnabled(True)
        self._planned = True
        try:
            data = json.loads(message)
            ok = data['ok']
            total = data['total']
            details = data['details']

            self.progress.setMaximum(total)
            self.progress.setValue(ok)
            self.progress.setFormat(f'Reachable {ok}/{total}')

            self._vp_reachable = [False] * len(self.viewpoints)
            for d in details:
                idx = d['index']
                reachable = d['reachable']
                self._vp_reachable[idx] = reachable
                if reachable:
                    self._set_vp_status(idx, 'Reachable', '#4CAF50')
                else:
                    self._set_vp_status(idx, 'Unreachable', '#F44336')

            self._log(f'Plan: {ok}/{total} viewpoints reachable')
            self.btn_exec.setEnabled(False)  # enable after selecting a VP
        except (json.JSONDecodeError, KeyError):
            self.progress.setFormat(message[:40])
            self._log(f'Plan result: {message}')
            self.btn_exec.setEnabled('Planned' in message or 'Computed' in message)

    def _on_exec_result(self, message: str):
        self.btn_plan.setEnabled(True)
        try:
            data = json.loads(message)
            idx = data['index']
            success = data['success']
            msg = data['message']
            if success:
                self._set_vp_status(idx, 'Executed', '#2196F3')
            else:
                self._set_vp_status(idx, 'Failed', '#F44336')
            self.progress.setFormat(msg)
            self._log(msg)
        except (json.JSONDecodeError, KeyError):
            self.progress.setFormat(message[:40])
            self._log(f'Exec result: {message}')
        self._on_selection_changed()

    def _on_targets(self, count: int):
        self._log(f'Received {count} camera target poses')

    def _on_selection_changed(self):
        if not self._planned:
            return
        rows = self.table.selectionModel().selectedRows()
        if not rows:
            self.btn_exec.setEnabled(False)
            return
        row = rows[0].row()
        self.btn_exec.setEnabled(self._vp_reachable[row])

    def _set_vp_status(self, row, text, color):
        item = self.table.item(row, 3)
        if item:
            item.setText(text)
            item.setForeground(QColor(color))

    def _reset_table_status(self):
        for row in range(self.table.rowCount()):
            item = self.table.item(row, 3)
            if item:
                item.setText('Pending')
                item.setForeground(QColor('#999'))

    def _log(self, text):
        self.log_text.append(text)


# --------------------------------------------------------------------------
# main
# --------------------------------------------------------------------------
def main(args=None):
    rclpy.init(args=args)
    bridge = RosBridge()

    node = DashboardNode(bridge)

    # Load viewpoints for table display
    import os
    from ament_index_python.packages import get_package_share_directory
    pkg_share = get_package_share_directory('visual_inspect')
    json_path = os.path.join(pkg_share, 'resource', 'rocket.json')
    _, viewpoints = load_viewpoints(json_path)

    # Spin ROS2 in a background thread
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    # Qt main loop
    app = QApplication(sys.argv)
    app.setStyle('Fusion')
    window = DashboardWindow(node, bridge, viewpoints)
    window.show()

    # Allow SIGINT / SIGTERM to close the Qt event loop
    def _shutdown_handler(*_args):
        window._pose_timer.stop()
        app.quit()
    signal.signal(signal.SIGINT, _shutdown_handler)
    signal.signal(signal.SIGTERM, _shutdown_handler)
    # Timer to let Python process signals inside Qt loop
    _sig_timer = QTimer()
    _sig_timer.timeout.connect(lambda: None)
    _sig_timer.start(200)

    exit_code = app.exec_()

    executor.shutdown()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(exit_code)

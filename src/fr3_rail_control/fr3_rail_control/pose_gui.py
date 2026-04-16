#!/usr/bin/env python3
"""
pose_gui.py
===========
Interface Qt5 pour envoyer manuellement une pose cible au mission_coordinator.
Publie sur /fr3_rail/target_pose (geometry_msgs/PoseStamped, frame world).

Lancer avec :
    ros2 run fr3_rail_control pose_gui
"""

import sys
import math
import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String

from PyQt5.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QDoubleSpinBox, QPushButton, QGroupBox, QTextEdit,
)
from PyQt5.QtCore import Qt, pyqtSignal, QObject


# ── Helper : quaternion depuis RPY (sans dépendance tf_transformations) ──────

def rpy_to_quaternion(roll, pitch, yaw):
    cr, sr = math.cos(roll * 0.5),  math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5),   math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,   # x
        cr * sp * cy + sr * cp * sy,   # y
        cr * cp * sy - sr * sp * cy,   # z
        cr * cp * cy + sr * sp * sy,   # w
    )


# ── Bridge pour émettre des signaux Qt depuis le thread ROS ──────────────────

class RosBridge(QObject):
    status_received = pyqtSignal(str)


# ── Widget principal ──────────────────────────────────────────────────────────

class PoseWidget(QWidget):

    def __init__(self, node: Node, bridge: RosBridge):
        super().__init__()
        self._node   = node
        self._bridge = bridge
        self._pub    = node.create_publisher(PoseStamped, '/fr3_rail/target_pose', 1)

        bridge.status_received.connect(self._append_status)

        self.setWindowTitle('PercuCob — Pose GUI')
        self._build_ui()

    # ── UI ────────────────────────────────────────────────────────────────────

    def _build_ui(self):
        root = QVBoxLayout()

        # Position XYZ
        pos_box = QGroupBox('Position cible (m, frame world)')
        pl = QHBoxLayout()
        self._x = self._labeled_spin('X', -1.0,  1.0,  0.0)
        self._y = self._labeled_spin('Y', -1.0,  2.0,  0.5)
        self._z = self._labeled_spin('Z',  0.0,  2.0,  1.1)
        for w in (self._x, self._y, self._z):
            pl.addWidget(w)
        pos_box.setLayout(pl)
        root.addWidget(pos_box)

        # Orientation RPY
        ori_box = QGroupBox('Orientation (deg, RPY)')
        ol = QHBoxLayout()
        self._roll  = self._labeled_spin('Roll',  -180, 180,   0)
        self._pitch = self._labeled_spin('Pitch', -180, 180, 180)   # Z vers patient
        self._yaw   = self._labeled_spin('Yaw',   -180, 180,   0)
        for w in (self._roll, self._pitch, self._yaw):
            ol.addWidget(w)
        ori_box.setLayout(ol)
        root.addWidget(ori_box)

        # Bouton envoi
        btn = QPushButton('Envoyer la pose')
        btn.setStyleSheet(
            'background-color:#1976D2; color:white; font-size:14px; padding:8px;')
        btn.clicked.connect(self._send_pose)
        root.addWidget(btn)

        # Log status
        root.addWidget(QLabel('Status :'))
        self._log = QTextEdit()
        self._log.setReadOnly(True)
        self._log.setMaximumHeight(130)
        root.addWidget(self._log)

        self.setLayout(root)
        self.resize(500, 400)

    def _labeled_spin(self, label, lo, hi, default) -> QGroupBox:
        box = QGroupBox(label)
        box.setAlignment(Qt.AlignCenter)
        inner = QVBoxLayout()
        sb = QDoubleSpinBox()
        sb.setRange(lo, hi)
        sb.setValue(default)
        sb.setSingleStep(0.01)
        sb.setDecimals(3)
        inner.addWidget(sb)
        box.setLayout(inner)
        return box

    @staticmethod
    def _val(group_box: QGroupBox) -> float:
        return group_box.findChild(QDoubleSpinBox).value()

    # ── Actions ───────────────────────────────────────────────────────────────

    def _send_pose(self):
        r = math.radians(self._val(self._roll))
        p = math.radians(self._val(self._pitch))
        y = math.radians(self._val(self._yaw))
        qx, qy, qz, qw = rpy_to_quaternion(r, p, y)

        msg = PoseStamped()
        msg.header.stamp    = self._node.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        msg.pose.position.x = self._val(self._x)
        msg.pose.position.y = self._val(self._y)
        msg.pose.position.z = self._val(self._z)
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw

        self._pub.publish(msg)
        self._append_status(
            f'Pose envoyee : ({msg.pose.position.x:.3f}, '
            f'{msg.pose.position.y:.3f}, {msg.pose.position.z:.3f})')

    def _append_status(self, text: str):
        self._log.append(text)


# ── Main ──────────────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node('pose_gui_node')

    bridge = RosBridge()

    # Abonnement au topic status depuis le noeud ROS
    node.create_subscription(
        String, '/fr3_rail/status',
        lambda msg: bridge.status_received.emit(msg.data),
        10)

    app = QApplication(sys.argv)
    gui = PoseWidget(node, bridge)
    gui.show()

    # Thread ROS en arrière-plan
    ros_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    ret = app.exec_()
    rclpy.shutdown()
    sys.exit(ret)


if __name__ == '__main__':
    main()

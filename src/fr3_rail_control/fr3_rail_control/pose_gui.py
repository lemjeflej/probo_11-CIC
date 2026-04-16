#!/usr/bin/env python3
"""
pose_gui.py
===========
Interface Qt5 pour envoyer une pose cible au cic_commander.
Publie sur /fr3_rail/target_pose (PoseStamped, frame world).
Affiche la pose TCP courante via TF2 et les limites de l'espace de travail.
"""

import signal
import sys
import math
import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String

import tf2_ros
from tf2_ros import Buffer, TransformListener

from PyQt5.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QLabel, QDoubleSpinBox, QPushButton, QGroupBox, QTextEdit,
)
from PyQt5.QtCore import Qt, pyqtSignal, QObject, QTimer
from PyQt5.QtGui import QFont


# ── Conversions RPY ↔ quaternion ──────────────────────────────────────────────

def quaternion_to_rpy(qx, qy, qz, qw):
    """Retourne (roll, pitch, yaw) en radians (convention ZYX)."""
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
    pitch = math.asin(sinp)
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def rpy_to_quaternion(roll, pitch, yaw):
    cr, sr = math.cos(roll * 0.5),  math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5),   math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


# ── Limites espace de travail (frame world) ───────────────────────────────────
# fr3_link0 à y = -0.85 + rail_pos dans world, reach max ≈ 0.70 m
# X et Z sont fixes ; Y se translate avec rail_pos.
WS_X = (-0.70,  0.70)
WS_Y_BASE = (-1.55, -0.10)   # pour rail_pos = 0
WS_Z = ( 0.35,  1.75)

# ── Positions des sphères cibles (frame world) ────────────────────────────────
# Cylindre patient à x=0.52, r_cylindre=0.12 → face robot à x=0.40
# Sphère tangente : centre à x = 0.40 - r_sphere = 0.38
SPHERES = [
    (0.38, 0.58, 1.12),   # Sphère 1 – côté robot, haut
    (0.52, 0.40, 1.26),   # Sphère 2 – haut du cylindre (sommet Z)
    (0.38, 0.25, 1.12),   # Sphère 3 – côté robot, bas-milieu
]

def ws_limits(rail_pos: float):
    """Retourne les limites workspace en world frame pour une position rail donnée."""
    return {
        'X': WS_X,
        'Y': (WS_Y_BASE[0] + rail_pos, WS_Y_BASE[1] + rail_pos),
        'Z': WS_Z,
    }


# ── Bridge Qt ↔ thread ROS ────────────────────────────────────────────────────

class RosBridge(QObject):
    status_received  = pyqtSignal(str)
    tcp_pose_updated = pyqtSignal(float, float, float, float, float, float, float)
    rail_pos_updated = pyqtSignal(float)


# ── Widget principal ──────────────────────────────────────────────────────────

class PoseWidget(QWidget):

    def __init__(self, node: Node, bridge: RosBridge):
        super().__init__()
        self._node   = node
        self._bridge = bridge
        self._mission_pub = node.create_publisher(PoseStamped, '/fr3_rail/mission_request', 1)

        self._tf_buffer   = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, node)

        self._rail_pos = 0.0   # position rail courante

        bridge.status_received.connect(self._append_status)
        bridge.tcp_pose_updated.connect(self._refresh_tcp)
        bridge.rail_pos_updated.connect(self._refresh_rail)

        self.setWindowTitle('PercuCob — Pose GUI')
        self._build_ui()

        self._tf_timer = QTimer(self)
        self._tf_timer.timeout.connect(self._poll_tf)
        self._tf_timer.start(100)   # 10 Hz

    # ── Construction UI ───────────────────────────────────────────────────────

    def _build_ui(self):
        root = QVBoxLayout()
        root.setSpacing(6)

        # Pose TCP courante
        tcp_box = QGroupBox('Pose TCP courante (frame world)')
        tl = QGridLayout()
        tl.setHorizontalSpacing(12)
        mono = QFont('Monospace')
        mono.setStyleHint(QFont.TypeWriter)

        def val_lbl():
            l = QLabel('---')
            l.setFont(mono)
            l.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            return l

        tl.addWidget(QLabel('X (m):'),    0, 0); self._lx = val_lbl(); tl.addWidget(self._lx, 0, 1)
        tl.addWidget(QLabel('Y (m):'),    0, 2); self._ly = val_lbl(); tl.addWidget(self._ly, 0, 3)
        tl.addWidget(QLabel('Z (m):'),    0, 4); self._lz = val_lbl(); tl.addWidget(self._lz, 0, 5)
        tl.addWidget(QLabel('Roll (°):'), 1, 0); self._lr = val_lbl(); tl.addWidget(self._lr, 1, 1)
        tl.addWidget(QLabel('Pitch (°):'),1, 2); self._lp = val_lbl(); tl.addWidget(self._lp, 1, 3)
        tl.addWidget(QLabel('Yaw (°):'),  1, 4); self._lyw = val_lbl(); tl.addWidget(self._lyw, 1, 5)
        tcp_box.setLayout(tl)
        root.addWidget(tcp_box)

        # Limites workspace (dynamiques selon position rail)
        self._ws_box = QGroupBox('Limites espace de travail  |  Rail : 0.00 m')
        wl = QHBoxLayout()
        self._ws_labels = {}
        for axis in ('X', 'Y', 'Z'):
            lo, hi = ws_limits(0.0)[axis]
            lbl = QLabel(f'<b>{axis}</b> : {lo:+.2f} → {hi:+.2f} m')
            lbl.setAlignment(Qt.AlignCenter)
            wl.addWidget(lbl)
            self._ws_labels[axis] = lbl
        self._ws_box.setLayout(wl)
        root.addWidget(self._ws_box)

        # Position cible
        pos_box = QGroupBox('Position cible (m, frame world)')
        pl = QHBoxLayout()
        self._x = self._spin('X', -1.0,  1.0,  0.0)
        self._y = self._spin('Y', -1.6,  0.0, -0.85)
        self._z = self._spin('Z',  0.3,  1.8,  1.2)
        for w in (self._x, self._y, self._z):
            pl.addWidget(w)
        pos_box.setLayout(pl)
        root.addWidget(pos_box)

        # Orientation RPY
        ori_box = QGroupBox('Orientation (deg, RPY)')
        ol = QHBoxLayout()
        self._roll  = self._spin('Roll',  -180, 180,   0)
        self._pitch = self._spin('Pitch', -180, 180, 180)
        self._yaw   = self._spin('Yaw',   -180, 180,   0)
        for w in (self._roll, self._pitch, self._yaw):
            ol.addWidget(w)
        ori_box.setLayout(ol)
        root.addWidget(ori_box)

        # Bouton unique : déplacement rail optimal + bras
        btn_send = QPushButton('Envoyer')
        btn_send.setStyleSheet(
            'background-color:#1976D2; color:white; font-size:14px; padding:10px;')
        btn_send.setToolTip(
            'Calcule la position rail optimale via la carte de capacité,\n'
            'déplace le rail, puis envoie la pose au CIC.')
        btn_send.clicked.connect(self._send_mission)
        root.addWidget(btn_send)

        # Sphères cibles
        sphere_box = QGroupBox('Cibles sphères')
        sl = QHBoxLayout()
        for i, (sx, sy, sz) in enumerate(SPHERES):
            btn = QPushButton(f'Sphère {i + 1}')
            btn.setStyleSheet(
                'background-color:#b71c1c; color:white; font-size:12px; padding:8px;')
            btn.setToolTip(f'TCP → ({sx:.2f}, {sy:.2f}, {sz:.2f}) m')
            btn.clicked.connect(lambda checked, idx=i: self._goto_sphere(idx))
            sl.addWidget(btn)
        sphere_box.setLayout(sl)
        root.addWidget(sphere_box)

        # Log
        root.addWidget(QLabel('Status :'))
        self._log = QTextEdit()
        self._log.setReadOnly(True)
        self._log.setMaximumHeight(100)
        root.addWidget(self._log)

        self.setLayout(root)
        self.resize(560, 520)

    def _spin(self, label, lo, hi, default) -> QGroupBox:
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
    def _val(gb: QGroupBox) -> float:
        return gb.findChild(QDoubleSpinBox).value()

    # ── Lecture TF2 ───────────────────────────────────────────────────────────

    def _poll_tf(self):
        try:
            t = self._tf_buffer.lookup_transform(
                'world', 'sonde_tcp', rclpy.time.Time())
            tr = t.transform.translation
            ro = t.transform.rotation
            self._bridge.tcp_pose_updated.emit(
                tr.x, tr.y, tr.z, ro.x, ro.y, ro.z, ro.w)
        except (tf2_ros.LookupException,
                tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException):
            pass

    def _refresh_tcp(self, tx, ty, tz, qx, qy, qz, qw):
        roll, pitch, yaw = quaternion_to_rpy(qx, qy, qz, qw)
        self._lx.setText(f'{tx:+.4f}')
        self._ly.setText(f'{ty:+.4f}')
        self._lz.setText(f'{tz:+.4f}')
        self._lr.setText(f'{math.degrees(roll):+.1f}°')
        self._lp.setText(f'{math.degrees(pitch):+.1f}°')
        self._lyw.setText(f'{math.degrees(yaw):+.1f}°')

        ws = ws_limits(self._rail_pos)
        for lbl, axis, val in [(self._lx, 'X', tx), (self._ly, 'Y', ty), (self._lz, 'Z', tz)]:
            lo, hi = ws[axis]
            lbl.setStyleSheet(f'color: {"#c62828" if val < lo or val > hi else "#1b5e20"};')

    def _refresh_rail(self, rail_pos: float):
        self._rail_pos = rail_pos
        ws = ws_limits(rail_pos)
        self._ws_box.setTitle(f'Limites espace de travail  |  Rail : {rail_pos:.3f} m')
        for axis, (lo, hi) in ws.items():
            self._ws_labels[axis].setText(f'<b>{axis}</b> : {lo:+.2f} → {hi:+.2f} m')

    # ── Envoi pose ────────────────────────────────────────────────────────────

    def _goto_sphere(self, idx: int):
        """Envoie le TCP au centre de la sphère idx (0-2) via mission coordinator."""
        sx, sy, sz = SPHERES[idx]
        r = math.radians(self._val(self._roll))
        p = math.radians(self._val(self._pitch))
        y = math.radians(self._val(self._yaw))
        qx, qy, qz, qw = rpy_to_quaternion(r, p, y)

        msg = PoseStamped()
        msg.header.stamp    = self._node.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        msg.pose.position.x = sx
        msg.pose.position.y = sy
        msg.pose.position.z = sz
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw

        self._mission_pub.publish(msg)
        self._append_status(
            f'[Sphère {idx + 1}] ({sx:.2f}, {sy:.2f}, {sz:.2f}) → mission coordinator')

    def _send_mission(self):
        """Publie sur /fr3_rail/mission_request → cic_mission_coordinator orchestre."""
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

        self._mission_pub.publish(msg)
        self._append_status(
            f'[Mission] Requete : ({msg.pose.position.x:.3f}, '
            f'{msg.pose.position.y:.3f}, {msg.pose.position.z:.3f}) '
            f'→ cic_mission_coordinator')

    def _append_status(self, text: str):
        self._log.append(text)


# ── Main ──────────────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node('pose_gui_node')

    bridge = RosBridge()
    node.create_subscription(
        String, '/fr3_rail/status',
        lambda msg: bridge.status_received.emit(msg.data), 10)

    def _on_joint_state(msg: JointState):
        if 'rail_joint' in msg.name:
            idx = msg.name.index('rail_joint')
            if idx < len(msg.position):
                bridge.rail_pos_updated.emit(msg.position[idx])

    node.create_subscription(JointState, '/joint_states', _on_joint_state, 10)

    app = QApplication(sys.argv)
    signal.signal(signal.SIGINT, lambda *_: app.quit())

    gui = PoseWidget(node, bridge)
    gui.show()

    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    ret = app.exec_()
    rclpy.shutdown()
    sys.exit(ret)


if __name__ == '__main__':
    main()

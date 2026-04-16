#!/usr/bin/env python3
"""
cic_mission_coordinator.py
==========================
Orchestre la stratégie de placement optimal du rail + suivi CIC :

  1. Reçoit une cible (x, y, z, roll, pitch, yaw) via /fr3_rail/mission_request
  2. Charge la carte de capacité (fr3_rail_carte)
  3. Calcule la position rail optimale (manipulabilité max)
  4. Commande le rail_controller (FollowJointTrajectory) → rail en position
  5. Met à jour le paramètre rail_position de cic_commander
  6. Publie la pose cible sur /fr3_rail/target_pose → CIC prend le relais

Topics :
  /fr3_rail/mission_request  — geometry_msgs/PoseStamped  (entrée)
  /fr3_rail/target_pose      — geometry_msgs/PoseStamped  (sortie → cic_commander)
  /fr3_rail/status           — std_msgs/String            (feedback)

Action :
  /rail_controller/follow_joint_trajectory  — FollowJointTrajectory

Lancer :
  ros2 run fr3_rail_control cic_mission_coordinator
"""

import math
import pickle
import os
import threading
import time

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory
from builtin_interfaces.msg import Duration

try:
    from ament_index_python.packages import get_package_share_directory
    _CARTE_DIR = os.path.join(
        get_package_share_directory('fr3_rail_carte'), 'results')
except Exception:
    _CARTE_DIR = os.path.join(
        os.path.dirname(__file__), '..', '..', '..', '..', '..', '..', '..',
        'fr3_rail_carte', 'results')


# ── Géométrie (identique à cic_commander.cpp) ─────────────────────────────────
Y_OFFSET_BASE = -0.85
Z_OFFSET      =  1.04
RAIL_MIN, RAIL_MAX, RAIL_STEP = 0.0, 1.7, 0.05
Z_VALUES = [0.00, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30]

RAIL_TRAVEL_TIME = 5.0   # secondes allouées au déplacement du rail


def _load_map():
    all_data = []
    for z in Z_VALUES:
        path = os.path.join(_CARTE_DIR, f"voxels_Z_{z:.2f}.pkl")
        with open(path, "rb") as f:
            all_data.extend(pickle.load(f))
    vpos   = np.array([v["voxel"]     for v in all_data])
    manips = np.array([v["manip_avg"] for v in all_data])
    accs   = np.array([v["acc"]       for v in all_data])
    return vpos, manips, accs


def _world_to_robot(target_world, rail_pos):
    x, y, z = target_world
    return np.array([x, y - (Y_OFFSET_BASE + rail_pos), z - Z_OFFSET])


def _find_optimal_rail(target_world, vpos, manips, accs):
    best_rp, best_m = 0.0, -1.0
    for rp in np.arange(RAIL_MIN, RAIL_MAX + RAIL_STEP, RAIL_STEP):
        tr    = _world_to_robot(target_world, rp)
        dists = np.linalg.norm(vpos - tr, axis=1)
        idx   = np.argmin(dists)
        if manips[idx] > best_m:
            best_m, best_rp = manips[idx], rp
    return best_rp, best_m


class CicMissionCoordinator(Node):

    def __init__(self):
        super().__init__('cic_mission_coordinator')

        # Chargement carte
        try:
            self._vpos, self._manips, self._accs = _load_map()
            self.get_logger().info(
                f'Carte chargee : {len(self._vpos)} voxels')
        except Exception as e:
            self.get_logger().error(f'Impossible de charger la carte : {e}')
            self._vpos = None

        # Publisher cible bras
        self._pose_pub = self.create_publisher(
            PoseStamped, '/fr3_rail/target_pose', 1)

        # Publisher status
        self._status_pub = self.create_publisher(
            String, '/fr3_rail/status', 10)

        # Subscriber requête mission
        self._req_sub = self.create_subscription(
            PoseStamped, '/fr3_rail/mission_request',
            self._on_mission_request, 1)

        # Action client rail
        self._rail_ac = ActionClient(
            self, FollowJointTrajectory,
            '/rail_controller/follow_joint_trajectory')

        self._busy = False
        self.get_logger().info('cic_mission_coordinator pret.')
        self._pub_status('Mission coordinator pret — en attente de requete.')

    # ── Requête de mission ────────────────────────────────────────────────────

    def _on_mission_request(self, msg: PoseStamped):
        if self._busy:
            self._pub_status('Mission en cours, requete ignoree.')
            return
        threading.Thread(target=self._run_mission, args=(msg,), daemon=True).start()

    def _run_mission(self, msg: PoseStamped):
        self._busy = True
        p = msg.pose.position
        target_world = (p.x, p.y, p.z)
        self._pub_status(
            f'Mission : cible ({p.x:.3f}, {p.y:.3f}, {p.z:.3f})')

        # ── 1. Position rail optimale ────────────────────────────────────────
        if self._vpos is None:
            self._pub_status('ERREUR : carte non chargee.')
            self._busy = False
            return

        rail_opt, manip = _find_optimal_rail(
            target_world, self._vpos, self._manips, self._accs)
        self._pub_status(
            f'Rail optimal : {rail_opt:.2f} m  (manip={manip:.4f})')

        # ── 2. Déplacement rail ──────────────────────────────────────────────
        if not self._rail_ac.wait_for_server(timeout_sec=5.0):
            self._pub_status('ERREUR : rail_controller non disponible.')
            self._busy = False
            return

        goal = FollowJointTrajectory.Goal()
        traj = JointTrajectory()
        traj.joint_names = ['rail_joint']
        pt = JointTrajectoryPoint()
        pt.positions  = [rail_opt]
        pt.velocities = [0.0]
        secs = int(RAIL_TRAVEL_TIME)
        pt.time_from_start = Duration(sec=secs, nanosec=0)
        traj.points = [pt]
        goal.trajectory = traj

        self._pub_status(f'Deplacement rail → {rail_opt:.2f} m...')
        future = self._rail_ac.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)

        goal_handle = future.result()
        if goal_handle is None or not goal_handle.accepted:
            self._pub_status('ERREUR : goal rail refuse.')
            self._busy = False
            return

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(
            self, result_future, timeout_sec=RAIL_TRAVEL_TIME + 3.0)
        self._pub_status('Rail en position.')

        # ── 3. Attente courte pour que /joint_states reflète la position finale
        # cic_commander lit rail_pos depuis joint_states — pas de set_parameters nécessaire
        time.sleep(0.3)

        # ── 4. Envoi pose cible au CIC ───────────────────────────────────────
        self._pose_pub.publish(msg)
        self._pub_status(
            f'Pose envoyee au CIC : ({p.x:.3f}, {p.y:.3f}, {p.z:.3f})')

        self._busy = False

    def _pub_status(self, text: str):
        self.get_logger().info(text)
        self._status_pub.publish(String(data=text))


def main(args=None):
    rclpy.init(args=args)
    node = CicMissionCoordinator()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()

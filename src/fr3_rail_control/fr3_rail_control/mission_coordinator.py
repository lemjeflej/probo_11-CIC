#!/usr/bin/env python3
"""
mission_coordinator.py
======================
Orchestre une mission PercuCob :
  1. Reçoit une pose cible (frame world) via /fr3_rail/target_pose
  2. Cherche la position rail optimale (appel service IK sur N candidats)
  3. Déplace le rail puis le bras en séquence

Topics :
  /fr3_rail/target_pose  [geometry_msgs/PoseStamped]  <- entrée
  /fr3_rail/status       [std_msgs/String]             -> état courant

Services appelés :
  /cartesian_commander/ik_solve  (fr3_rail_control/srv/IKSolve)

Actions appelées :
  /rail_controller/follow_joint_trajectory
  /arm_controller/follow_joint_trajectory

À l'étape 5, _find_best_rail sera remplacée par optimal_rail_finder
qui lit la carte de capacité pour choisir la position rail optimale.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration

from fr3_rail_control.srv import IKSolve


ARM_JOINTS = [
    'fr3_joint1', 'fr3_joint2', 'fr3_joint3', 'fr3_joint4',
    'fr3_joint5', 'fr3_joint6', 'fr3_joint7',
]

# Positions rail candidates (m) — 16 points sur [0.1, 1.6]
# Remplacées à l'étape 5 par la carte de capacité
RAIL_CANDIDATES = [0.1 + i * (1.5 / 15) for i in range(16)]

MOVE_DURATION_SEC = 5


class MissionCoordinator(Node):

    def __init__(self):
        super().__init__('mission_coordinator')

        # Callback groups séparés pour éviter les deadlocks
        # (la subscription ne bloque pas les clients)
        self._sub_cbg  = MutuallyExclusiveCallbackGroup()
        self._cli_cbg  = MutuallyExclusiveCallbackGroup()

        # Service IK
        self._ik_client = self.create_client(
            IKSolve, '/cartesian_commander/ik_solve',
            callback_group=self._cli_cbg)

        # Action clients controllers
        self._rail_ac = ActionClient(
            self, FollowJointTrajectory,
            '/rail_controller/follow_joint_trajectory')
        self._arm_ac = ActionClient(
            self, FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory')

        # Topic status
        self._status_pub = self.create_publisher(String, '/fr3_rail/status', 10)

        # Entrée pose cible
        self._pose_sub = self.create_subscription(
            PoseStamped, '/fr3_rail/target_pose',
            self._on_target_pose, 1,
            callback_group=self._sub_cbg)

        self.get_logger().info('mission_coordinator pret.')

    # ── Entrée principale ─────────────────────────────────────────────────────

    def _on_target_pose(self, msg: PoseStamped):
        self._pub_status('Recherche IK...')

        result = self._find_best_rail(msg)
        if result is None:
            self._pub_status('Aucune solution IK sur toute la plage rail.')
            self.get_logger().error('IK echoue pour tous les candidats rail.')
            return

        rail_pos, joint_pos = result
        self.get_logger().info(f'Position rail optimale : {rail_pos:.3f} m')

        self._pub_status(f'Deplacement rail -> {rail_pos:.2f} m...')
        if not self._move_rail(rail_pos):
            self._pub_status('Erreur mouvement rail.')
            return

        self._pub_status('Deplacement bras...')
        if self._move_arm(joint_pos):
            self._pub_status(f'Cible atteinte (rail = {rail_pos:.2f} m).')
        else:
            self._pub_status('Erreur mouvement bras.')

    # ── Recherche de la position rail optimale ────────────────────────────────

    def _find_best_rail(self, pose_stamped: PoseStamped):
        """
        Itère sur RAIL_CANDIDATES, retourne (rail_pos, joint_positions)
        du premier candidat pour lequel l'IK converge.

        À l'étape 5, cette méthode sera remplacée par optimal_rail_finder
        qui maximise la manipulabilité sur la carte de capacité.
        """
        if not self._ik_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('Service /cartesian_commander/ik_solve non disponible.')
            return None

        for rail_pos in RAIL_CANDIDATES:
            req = IKSolve.Request()
            req.target_pose  = pose_stamped.pose
            req.rail_position = float(rail_pos)
            req.seed_positions = []   # utilise la posture home par défaut

            future = self._ik_client.call_async(req)
            rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)

            if future.result() is not None and future.result().success:
                self.get_logger().info(
                    f'IK OK pour rail={rail_pos:.3f} m  '
                    f'({future.result().message})')
                return float(rail_pos), list(future.result().joint_positions)

        return None

    # ── Mouvements ────────────────────────────────────────────────────────────

    def _move_rail(self, position: float) -> bool:
        return self._exec_trajectory(
            self._rail_ac, ['rail_joint'], [position], MOVE_DURATION_SEC, 'rail')

    def _move_arm(self, positions) -> bool:
        return self._exec_trajectory(
            self._arm_ac, ARM_JOINTS, positions, MOVE_DURATION_SEC, 'bras')

    def _exec_trajectory(self, ac, joint_names, positions, duration_sec, label) -> bool:
        ac.wait_for_server()

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = joint_names
        pt = JointTrajectoryPoint()
        pt.positions  = [float(p) for p in positions]
        pt.velocities = [0.0] * len(positions)
        pt.time_from_start = Duration(sec=duration_sec, nanosec=0)
        goal.trajectory.points = [pt]

        future = ac.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()

        if not handle.accepted:
            self.get_logger().error(f'[{label}] goal refuse')
            return False

        res_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_future)
        ok = res_future.result().status == 4   # GoalStatus.STATUS_SUCCEEDED
        self.get_logger().info(f'[{label}] {"succes" if ok else "echec"}')
        return ok

    # ── Utilitaires ───────────────────────────────────────────────────────────

    def _pub_status(self, text: str):
        msg = String()
        msg.data = text
        self._status_pub.publish(msg)
        self.get_logger().info(f'STATUS: {text}')


def main(args=None):
    rclpy.init(args=args)
    node = MissionCoordinator()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""
test_sequence.py
================
Valide le séquençage rail → bras en CLI.

Usage :
    ros2 run fr3_rail_bringup test_sequence
    ros2 run fr3_rail_bringup test_sequence --ros-args -p rail_pos:=0.8
"""

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration


ARM_HOME = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
ARM_EXTENDED = [0.0, -0.3, 0.0, -1.5, 0.0, 1.2, 0.785]


class SequenceTest(Node):
    def __init__(self):
        super().__init__('sequence_test')

        self.declare_parameter('rail_pos', 0.6)
        self._rail_pos = self.get_parameter('rail_pos').value

        self._rail_client = ActionClient(
            self, FollowJointTrajectory,
            '/rail_controller/follow_joint_trajectory'
        )
        self._arm_client = ActionClient(
            self, FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory'
        )

    # ── helpers ──────────────────────────────────────────────────────────────

    def _make_goal(self, joint_names, positions, duration_sec):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = joint_names
        pt = JointTrajectoryPoint()
        pt.positions = [float(p) for p in positions]
        pt.velocities = [0.0] * len(positions)
        pt.time_from_start = Duration(sec=duration_sec, nanosec=0)
        goal.trajectory.points = [pt]
        return goal

    def _send_and_wait(self, client, goal, label):
        self.get_logger().info(f'[{label}] attente du serveur…')
        client.wait_for_server()
        self.get_logger().info(f'[{label}] envoi de la trajectoire…')
        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f'[{label}] goal refusé !')
            return False

        self.get_logger().info(f'[{label}] goal accepté, attente du résultat…')
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        result = result_future.result().result
        code = result_future.result().status
        # GoalStatus.STATUS_SUCCEEDED == 4
        if code == 4:
            self.get_logger().info(f'[{label}] succès ✓')
            return True
        else:
            self.get_logger().warn(f'[{label}] status={code}  error_code={result.error_code}')
            return False

    # ── séquence principale ───────────────────────────────────────────────────

    def run(self):
        # 1. Rail → rail_pos
        rail_goal = self._make_goal(
            ['rail_joint'], [self._rail_pos], duration_sec=5
        )
        ok = self._send_and_wait(self._rail_client, rail_goal, 'rail')
        if not ok:
            self.get_logger().error('Arrêt après échec rail.')
            return

        # 2. Bras → posture étendue
        arm_goal = self._make_goal(
            ['fr3_joint1', 'fr3_joint2', 'fr3_joint3',
             'fr3_joint4', 'fr3_joint5', 'fr3_joint6', 'fr3_joint7'],
            ARM_EXTENDED, duration_sec=5
        )
        self._send_and_wait(self._arm_client, arm_goal, 'bras')


def main(args=None):
    rclpy.init(args=args)
    node = SequenceTest()
    node.run()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

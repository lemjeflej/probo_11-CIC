"""
display.launch.py
=================
Visualisation URDF dans RViz — sans Gazebo, sans controllers.

Lance :
  - robot_state_publisher  (publie /robot_description + TF statique)
  - joint_state_publisher_gui  (sliders pour bouger les joints manuellement)
  - rviz2

Objectif étape 1 :
  Valider que l'arbre cinématique est correct :
    world → rail_base → [rail_joint] → rail_carriage → fr3_link0
    → fr3_joint1…7 → sonde_base → sonde_tcp

Usage :
  ros2 launch fr3_rail_bringup display.launch.py
"""

import os
import xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    desc_pkg   = get_package_share_directory('fr3_rail_description')
    bringup_pkg = get_package_share_directory('fr3_rail_bringup')

    # ── Traitement du xacro ──────────────────────────────────────────
    xacro_file = os.path.join(desc_pkg, 'urdf', 'fr3_rail.urdf.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    # ── RViz config ──────────────────────────────────────────────────
    rviz_config = os.path.join(bringup_pkg, 'config', 'fr3_rail.rviz')

    # ── Nœuds ────────────────────────────────────────────────────────
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='screen',
    )

    joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
    )

    return LaunchDescription([
        robot_state_publisher,
        joint_state_publisher_gui,
        rviz,
    ])
